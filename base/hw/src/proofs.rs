//! Kani bounded proofs for the pure building blocks.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`). Each harness states a
//! property over *all* inputs of the given bit width, so where a proptest
//! samples, these exhaust.

#![allow(dead_code)]

use core::time::Duration;

use crate::array_mmio::ArrayMmio;
use crate::bits::{Bits, Field, Register};
use crate::dma::{BusAddr, HostDma, Segment};
use crate::hal::NopHal;
use crate::mmio::{Mmio, Reg};
use crate::portio::{PortIo, PortWindow};
use crate::ring::{DescRing, DynShift, PhaseRing, Ring, Slot, WordRing};

/// Any `width` low bits mask has exactly `width` ones, for every width.
#[kani::proof]
fn low_mask_popcount() {
    let width: u32 = kani::any();
    kani::assume(width <= 32);
    let m = <u32 as Bits>::low_mask(width);
    assert_eq!(m.count_ones(), width);
}

/// `with` then `get` returns the value truncated to the field, and leaves
/// every other bit of the register untouched. Exhaustive over all 32-bit
/// registers, values, and field geometries.
#[kani::proof]
fn field_with_get_roundtrip_u32() {
    let shift: u32 = kani::any();
    let width: u32 = kani::any();
    kani::assume(width >= 1 && width <= 32 && shift < 32 && shift + width <= 32);
    let f: Field<u32> = Field::new(shift, width);
    let raw: u32 = kani::any();
    let v: u32 = kani::any();
    let out = raw.with(f, v);
    assert_eq!(out.get(f), v & f.max());
    assert_eq!(out & !f.mask(), raw & !f.mask());
    assert_eq!(out.without(f) & f.mask(), 0);
}

/// Same property for 64-bit registers.
#[kani::proof]
fn field_with_get_roundtrip_u64() {
    let shift: u32 = kani::any();
    let width: u32 = kani::any();
    kani::assume(width >= 1 && width <= 64 && shift < 64 && shift + width <= 64);
    let f: Field<u64> = Field::new(shift, width);
    let raw: u64 = kani::any();
    let v: u64 = kani::any();
    let out = raw.with(f, v);
    assert_eq!(out.get(f), v & f.max());
    assert_eq!(out & !f.mask(), raw & !f.mask());
}

/// Ring indices stay in range, `len + free == size - 1`, and push/pop
/// preserve the FIFO invariant for any reachable state.
#[kani::proof]
#[kani::unwind(4)]
fn ring_invariants() {
    let size: u32 = kani::any();
    kani::assume(size >= 2 && size <= 1 << 16);
    let head: u32 = kani::any();
    let tail: u32 = kani::any();
    kani::assume(head < size && tail < size);
    // Any (head, tail) pair with both in range is a reachable state.
    let mut r = Ring::new(size);
    assert!(r.set_head(head));
    assert!(r.set_tail(tail));
    let len = r.len();
    assert!(len < size);
    assert_eq!(len + r.free(), size - 1);
    assert_eq!(r.is_empty(), len == 0);
    assert_eq!(r.is_full(), len == size - 1);

    let op: u8 = kani::any();
    if op & 1 == 0 {
        let pushed = r.push();
        assert_eq!(pushed.is_some(), len < size - 1);
        if pushed.is_some() {
            assert_eq!(r.len(), len + 1);
            assert_eq!(pushed.unwrap().0, tail);
        }
    } else {
        let popped = r.pop();
        assert_eq!(popped.is_some(), len > 0);
        if popped.is_some() {
            assert_eq!(r.len(), len - 1);
            assert_eq!(popped.unwrap().0, head);
        }
    }
    assert!(r.head().0 < size && r.tail().0 < size);
}

/// Out-of-range head/tail from the device are rejected and leave the ring
/// unchanged.
#[kani::proof]
fn ring_rejects_bad_device_index() {
    let size: u32 = kani::any();
    kani::assume(size >= 2);
    let mut r = Ring::new(size);
    let before = r;
    let h: u32 = kani::any();
    kani::assume(h >= size);
    assert!(!r.set_head(h));
    assert!(!r.set_tail(h));
    assert_eq!(r, before);
}

/// `PhaseRing::advance` returns the slot it consumed, wraps to zero exactly
/// at `size`, and flips phase exactly then. One step from the initial state
/// and one step from the state just before wrap cover both branches; the
/// proptest in `ring.rs` covers arbitrary depth.
#[kani::proof]
#[kani::unwind(6)]
fn phase_ring_advance() {
    let size: u32 = kani::any();
    kani::assume(size >= 2 && size <= 3);
    let phase: bool = kani::any();
    let mut p = PhaseRing::new(size, phase);
    let mut expected_head = 0u32;
    let mut expected_phase = phase;
    let mut i = 0;
    while i < size + 1 {
        assert_eq!(p.head().0, expected_head);
        assert_eq!(p.expected_phase(), expected_phase);
        let s = p.advance();
        assert_eq!(s.0, expected_head);
        expected_head += 1;
        if expected_head == size {
            expected_head = 0;
            expected_phase = !expected_phase;
        }
        i += 1;
    }
}

crate::flags! {
    struct ProofFlags(u64) {
        A = 0, "A";
        B = 7, "B";
        C = 63, "C";
    }
}

/// `flags!` set algebra: `with` adds exactly the member's bit, `without`
/// removes exactly it, `contains`/`intersects` agree with the bit tests,
/// for every starting set.
#[kani::proof]
fn flags_set_algebra() {
    let raw: u64 = kani::any();
    let s = ProofFlags(raw);
    let members = [ProofFlags::A, ProofFlags::B, ProofFlags::C];
    let which: u8 = kani::any();
    kani::assume(which < 3);
    let m = members[which as usize];
    assert_eq!(s.with(m).0, raw | m.0);
    assert_eq!(s.without(m).0, raw & !m.0);
    assert!(s.with(m).contains(m));
    assert!(!s.without(m).contains(m));
    assert_eq!(s.contains(m), raw & m.0 != 0);
    assert_eq!(s.intersects(m), raw & m.0 != 0);
    assert!(s.contains(ProofFlags::NONE));
    assert_eq!(s.is_empty(), raw == 0);
    assert_eq!((s | m).0, s.with(m).0);
}

/// `DescRing` puts entry `i` at `i << shift`, owes a doorbell exactly
/// after a claim and never after a store, and the store carries the tail,
/// for every small geometry and every reachable claim count. One proof for
/// each size from two to four, with loops over all shifts and counts.
#[kani::proof]
#[kani::unwind(6)]
fn desc_ring_of_two() {
    desc_ring_offsets_and_doorbell(2);
}

#[kani::proof]
#[kani::unwind(6)]
fn desc_ring_of_three() {
    desc_ring_offsets_and_doorbell(3);
}

#[kani::proof]
#[kani::unwind(6)]
fn desc_ring_of_four() {
    desc_ring_offsets_and_doorbell(4);
}

fn desc_ring_offsets_and_doorbell(size: u32) {
    for shift in 0..=2 {
        for n in 0..=4 {
            desc_ring_claims(size, shift, n);
        }
    }
}

fn desc_ring_claims(size: u32, shift: u8, n: u32) {
    // 4 entries of at most 4 bytes.
    let mut r = DescRing::new(
        HostDma::new([0u8; 16], BusAddr(0x100)),
        size,
        DynShift(shift),
        1,
    )
    .unwrap();
    let hal = NopHal::new();
    let mmio = ArrayMmio::<1>::new();
    let db = Reg::<u32>::new(0);
    let mut i = 0;
    while i < n {
        let got = r.push(&[0xa5]);
        if i < size - 1 {
            let slot = got.unwrap();
            assert_eq!(slot.0, i);
            assert_eq!(r.offset(slot), (i as usize) << shift);
            assert_eq!(r.addr_of(slot).0, 0x100 + ((i as u64) << shift));
            assert_eq!(r.buffer().bytes()[(i as usize) << shift], 0xa5);
            assert!(r.needs_doorbell());
        } else {
            assert!(got.is_none());
        }
        i += 1;
    }
    let tail = r.ring_doorbell(&hal, &mmio, db);
    assert_eq!(tail, r.tail().0);
    assert_eq!(mmio.word(0), tail);
    assert!(!r.needs_doorbell());
    assert_eq!(r.rung_tail(), Slot(tail));
    assert_eq!(r.len() + r.free(), size - 1);
    // A poll-kick doorbell publishes the same tail and clears the debt.
    let pushed = r.push(&[1]).is_some();
    assert_eq!(r.needs_doorbell(), pushed);
    let t2 = r.ring_doorbell_with(&hal, || mmio.set_word(0, 0x40));
    assert_eq!(t2, r.tail().0);
    assert_eq!(mmio.word(0), 0x40);
    assert!(!r.needs_doorbell());
}

/// `Segment::end` is start plus length for every address and length that
/// fit, and `Register::is_all_ones` is exactly the all-ones test at every
/// width.
#[kani::proof]
fn segment_and_register_basics() {
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    kani::assume(addr <= u64::MAX - u64::from(u32::MAX));
    let s = Segment::new(BusAddr(addr), len);
    assert_eq!(s.end(), addr + u64::from(len));
    assert_eq!(s.is_empty(), len == 0);
    let a: u8 = kani::any();
    let b: u16 = kani::any();
    let c: u32 = kani::any();
    let d: u64 = kani::any();
    assert_eq!(a.is_all_ones(), a == u8::MAX);
    assert_eq!(b.is_all_ones(), b == u16::MAX);
    assert_eq!(c.is_all_ones(), c == u32::MAX);
    assert_eq!(d.is_all_ones(), d == u64::MAX);
    assert_eq!(ProofFlags(d).0, d);
}

/// `ByteSource` typed accessors over an array equal `from_le_bytes` of the
/// same bytes, for every byte pattern and every in-range offset.
#[kani::proof]
fn byte_source_accessors_are_little_endian() {
    use crate::bytes::ByteSource;
    let bytes: [u8; 16] = kani::any();
    let off: usize = kani::any();
    kani::assume(off <= 8);
    let s: &[u8] = &bytes;
    assert_eq!(
        s.u16_at(off),
        u16::from_le_bytes([bytes[off], bytes[off + 1]])
    );
    assert_eq!(
        bytes.u32_at(off),
        u32::from_le_bytes([bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]])
    );
    let mut w = [0u8; 8];
    w.copy_from_slice(&bytes[off..off + 8]);
    assert_eq!(s.u64_at(off), u64::from_le_bytes(w));
    assert_eq!(bytes.u8_at(off), bytes[off]);
    assert_eq!(
        s.array_at::<4>(off),
        [bytes[off], bytes[off + 1], bytes[off + 2], bytes[off + 3]]
    );
}

/// `PciConfig`'s narrow defaults land in exactly their bytes of the dword:
/// an 8- or 16-bit write followed by a read of the same offset returns the
/// value and leaves the other bytes of the dword untouched, for every
/// offset and every prior contents.
#[kani::proof]
fn pci_config_narrow_defaults() {
    use crate::pci::PciConfig;
    use core::cell::Cell;
    struct One(Cell<u32>);
    impl PciConfig for One {
        fn read32(&self, _: u16) -> u32 {
            self.0.get()
        }
        fn write32(&self, _: u16, v: u32) {
            self.0.set(v);
        }
    }
    let init: u32 = kani::any();
    let c = One(Cell::new(init));
    let off: u16 = kani::any();
    kani::assume(off < 4);
    let b: u8 = kani::any();
    c.write8(off, b);
    assert_eq!(c.read8(off), b);
    let shift = u32::from(off) * 8;
    assert_eq!(c.0.get() & !(0xff << shift), init & !(0xff << shift));
    let c = One(Cell::new(init));
    let off: u16 = kani::any();
    kani::assume(off == 0 || off == 2);
    let w: u16 = kani::any();
    c.write16(off, w);
    assert_eq!(c.read16(off), w);
    let shift = u32::from(off) * 8;
    assert_eq!(c.0.get() & !(0xffff << shift), init & !(0xffff << shift));
}

/// `PortWindow` maps byte offset `n` to port `base + n` at every width,
/// for every base and every offset that stays inside the 16-bit port
/// space, and forwards exactly the value written.
#[kani::proof]
fn port_window_offsets() {
    use core::cell::Cell;
    struct Last(Cell<(u16, u32, u8)>);
    impl PortIo for Last {
        fn inb(&self, port: u16) -> u8 {
            self.0.set((port, 0, 1));
            0x5a
        }
        fn outb(&self, port: u16, v: u8) {
            self.0.set((port, u32::from(v), 1));
        }
        fn inw(&self, port: u16) -> u16 {
            self.0.set((port, 0, 2));
            0x5a5a
        }
        fn outw(&self, port: u16, v: u16) {
            self.0.set((port, u32::from(v), 2));
        }
        fn inl(&self, port: u16) -> u32 {
            self.0.set((port, 0, 4));
            0x5a5a_5a5a
        }
        fn outl(&self, port: u16, v: u32) {
            self.0.set((port, v, 4));
        }
    }
    let base: u16 = kani::any();
    let offset: usize = kani::any();
    kani::assume(offset <= (u16::MAX - base) as usize);
    let io = Last(Cell::new((0, 0, 0)));
    let w = PortWindow::new(&io, base);
    let want = base + offset as u16;
    assert_eq!(w.port(offset), want);
    let b: u8 = kani::any();
    w.write8(offset, b);
    assert_eq!(io.0.get(), (want, u32::from(b), 1));
    assert_eq!(w.read8(offset), 0x5a);
    assert_eq!(io.0.get(), (want, 0, 1));
    let h: u16 = kani::any();
    w.write16(offset, h);
    assert_eq!(io.0.get(), (want, u32::from(h), 2));
    assert_eq!(w.read16(offset), 0x5a5a);
    let d: u32 = kani::any();
    w.write32(offset, d);
    assert_eq!(io.0.get(), (want, d, 4));
    assert_eq!(w.read32(offset), 0x5a5a_5a5a);
}

/// `ArrayMmio` as a configuration space: in-range dwords store and load
/// exactly, out-of-range reads are all ones and writes are dropped, for
/// every offset.
#[kani::proof]
fn array_mmio_config_space_bounds() {
    use crate::pci::PciConfig;
    let c = ArrayMmio::<4>::new();
    let off: u16 = kani::any();
    let v: u32 = kani::any();
    PciConfig::write32(&c, off, v);
    let r = PciConfig::read32(&c, off);
    if usize::from(off) < 16 {
        assert_eq!(r, v);
    } else {
        assert_eq!(r, u32::MAX);
        for i in 0..4 {
            assert_eq!(c.word(i * 4), 0);
        }
    }
}

/// `MsixCap` sizes: the table is 16 bytes per entry and the pending-bit
/// array holds one bit per entry in whole qwords, for every legal
/// `QSIZE` (1..=2048 entries).
#[kani::proof]
fn msix_cap_sizes() {
    let n: u16 = kani::any();
    kani::assume(n >= 1 && n <= 2048);
    let cap = crate::pci::MsixCap {
        offset: 0x40,
        table_size: n,
        table_bir: 0,
        table_offset: 0,
        pba_bir: 0,
        pba_offset: 0,
    };
    assert_eq!(cap.table_bytes(), usize::from(n) * 16);
    let pba = cap.pba_bytes();
    assert_eq!(pba % 8, 0);
    assert!(pba * 8 >= usize::from(n) && pba * 8 < usize::from(n) + 64);
}

/// `MsixTable`: a message written to any entry reads back, keeps the
/// entry's mask state, touches no other entry, and an out-of-range index
/// changes nothing.
#[kani::proof]
fn msix_table_write_read() {
    use crate::pci::{MsiMsg, MsixTable};
    let regs = ArrayMmio::<12>::new(); // three entries
    let t = MsixTable::new(&regs, 3);
    let masked: [bool; 3] = kani::any();
    for (i, m) in masked.iter().enumerate() {
        t.set_masked(i as u16, *m);
    }
    let idx: u16 = kani::any();
    let msg = MsiMsg {
        address: kani::any(),
        data: kani::any(),
    };
    let before: [u32; 12] = core::array::from_fn(|i| regs.word(i * 4));
    let ok = t.write_message(idx, msg);
    assert_eq!(ok, idx < 3);
    if ok {
        assert_eq!(t.read_message(idx), Some(msg));
        assert_eq!(t.is_masked(idx), masked[usize::from(idx)]);
        for w in 0..12 {
            if w / 4 != usize::from(idx) {
                assert_eq!(regs.word(w * 4), before[w]);
            }
        }
    } else {
        assert_eq!(t.read_message(idx), None);
        assert!(t.is_masked(idx));
        for w in 0..12 {
            assert_eq!(regs.word(w * 4), before[w]);
        }
    }
}

// ---------------------------------------------------------------------------
// Cohesion pass 4: TagSet, the extended-capability walk, Bound.
// ---------------------------------------------------------------------------

/// `reserve_in` takes exactly the lowest free tag inside `within`, or
/// reports `None` exactly when there is none, and keeps
/// `reserved ⊆ usable`. Exhaustive over every 32-bit state and mask.
#[kani::proof]
fn tagset_reserve_takes_the_lowest_free() {
    use crate::tags::TagSet;
    let usable: u32 = kani::any();
    let reserved: u32 = kani::any();
    let within: u32 = kani::any();
    let mut t = TagSet::from_raw(usable, reserved);
    let before = t.reserved();
    let free = usable & !before & within;
    match t.reserve_in(within) {
        None => {
            assert_eq!(free, 0);
            assert_eq!(t.reserved(), before);
        }
        Some(tag) => {
            assert_eq!(u32::from(tag), free.trailing_zeros());
            assert_eq!(t.reserved(), before | 1 << tag);
            assert_eq!(before & 1 << tag, 0);
        }
    }
    assert_eq!(t.reserved() & !t.usable(), 0);
}

/// `reserve_tag` succeeds exactly for a usable free tag; `release` clears
/// exactly that tag (any tag number, including ones past the mask).
#[kani::proof]
fn tagset_reserve_tag_and_release() {
    use crate::tags::TagSet;
    let usable: u32 = kani::any();
    let reserved: u32 = kani::any();
    let tag: u8 = kani::any();
    let mut t = TagSet::from_raw(usable, reserved);
    let before = t.reserved();
    let bit = if tag < 32 { 1u32 << tag } else { 0 };
    let ok = t.reserve_tag(tag);
    assert_eq!(ok, bit != 0 && usable & !before & bit != 0);
    assert_eq!(t.reserved(), if ok { before | bit } else { before });
    t.release(tag);
    assert_eq!(t.reserved(), before & !bit);
    assert_eq!(t.reserved() & !t.usable(), 0);
}

/// `drain(done)` yields exactly the reserved tags in `done`, each once,
/// lowest first, and leaves the rest reserved. Exhaustive over 8-bit sets.
#[kani::proof]
#[kani::unwind(10)]
fn tagset_drain_yields_done_and_reserved_in_order() {
    use crate::tags::TagSet;
    let usable: u8 = kani::any();
    let reserved: u8 = kani::any();
    let done: u8 = kani::any();
    let mut t = TagSet::from_raw(usable, reserved);
    let before = t.reserved();
    let mut seen: u8 = 0;
    let mut last: Option<u8> = None;
    let mut d = t.drain(done);
    assert_eq!(d.len(), (before & done).count_ones() as usize);
    while let Some(tag) = d.next() {
        assert!(tag < 8);
        assert!(last.is_none_or(|l| tag > l));
        assert_eq!(seen & 1 << tag, 0);
        seen |= 1 << tag;
        last = Some(tag);
    }
    assert_eq!(seen, before & done);
    assert_eq!(t.reserved(), before & !done);
}

/// The extended-capability walk reads at most `PCI_FIND_EXT_CAP_TTL` (480)
/// headers whatever the device returns, by induction over `next`:
///
/// * a walk starts with a budget of exactly 480 at `0x100`;
/// * from any state with offset dword aligned and below 4 KiB, one `next`
///   reads configuration space at most once, and either yields a
///   capability at that offset and spends exactly one unit of budget
///   (keeping the offset invariant for the next step), or ends the walk for
///   good (every later `next` is `None` and reads nothing).
///
/// So after 480 yields the budget is 0 and the walk is over. The device is
/// fully adversarial: every header read is arbitrary.
#[kani::proof]
fn ext_cap_walk_is_bounded() {
    use crate::pci::{ExtCapabilities, PCI_CFG_SPACE_SIZE, PCI_FIND_EXT_CAP_TTL, PciConfig};
    use core::cell::Cell;

    /// Configuration space that answers every read with something new.
    struct Adversary(Cell<u32>);
    impl PciConfig for Adversary {
        fn read32(&self, _: u16) -> u32 {
            self.0.set(self.0.get() + 1);
            kani::any()
        }
        fn write32(&self, _: u16, _: u32) {}
    }

    assert_eq!(PCI_FIND_EXT_CAP_TTL, 480);
    let cfg = Adversary(Cell::new(0));
    let fresh = ExtCapabilities::new(&cfg);
    assert_eq!(
        (fresh.pos(), fresh.ttl()),
        (PCI_CFG_SPACE_SIZE, PCI_FIND_EXT_CAP_TTL)
    );

    let pos: u16 = kani::any();
    let ttl: u16 = kani::any();
    kani::assume(pos < 4096 && pos % 4 == 0 && ttl <= PCI_FIND_EXT_CAP_TTL);
    let mut walk = ExtCapabilities::at(&cfg, pos, ttl);
    match walk.next() {
        Some(cap) => {
            assert!(ttl > 0);
            assert_eq!(walk.ttl(), ttl - 1);
            assert_eq!(cap.offset, pos);
            assert!(cap.offset >= PCI_CFG_SPACE_SIZE);
            assert!(walk.pos() < 4096 && walk.pos() % 4 == 0);
            assert_eq!(cfg.0.get(), 1);
        }
        None => {
            assert!(cfg.0.get() <= 1);
            let reads = cfg.0.get();
            assert!(walk.next().is_none());
            assert_eq!(cfg.0.get(), reads, "an ended walk reads nothing");
        }
    }
}

/// A bound's deadline is the start plus the limit, saturating at the end
/// of time, for every start and every limit (seconds up to 2^35, past the
/// 584 years a `u64` of nanoseconds holds, so both sides of saturation are
/// covered).
#[kani::proof]
#[kani::solver(kissat)]
fn bound_deadline_saturates() {
    use crate::time::Instant;
    use crate::wait::Bound;
    let start: u64 = kani::any();
    let secs: u64 = kani::any();
    let sub: u32 = kani::any();
    kani::assume(secs < 1 << 35 && sub < 1_000_000_000);
    let b = Bound::new(Duration::new(secs, sub), Duration::ZERO);
    let d = b.deadline(Instant::from_nanos(start));
    let limit = u128::from(secs) * 1_000_000_000 + u128::from(sub);
    let want = u128::from(start) + limit;
    let want = if want > u128::from(u64::MAX) {
        u64::MAX
    } else {
        want as u64
    };
    assert_eq!(d.as_nanos(), want);
    assert!(d >= Instant::from_nanos(start));
    assert_eq!(b.is_paced(), limit == 0);
    assert!(b.with_limit(Duration::ZERO).is_paced());
    assert_eq!(b.max_probes(), None);
    assert_eq!(b.with_limit(Duration::ZERO).poll, b.poll);
}

/// The wait loop (`wait::poll_until`'s shape) under a clock that advances
/// by at least `poll` per sleep probes at most `max_probes` times and
/// gives up no earlier than the limit.
///
/// By induction: the state before the first sleep is one of `reached`, a
/// sleep of any length leads from there to another one, and the loop ends
/// well from each. All of them are below `max_probes`, so the loop ends.
#[kani::proof]
fn bound_max_probes_covers_the_loop() {
    use crate::time::Instant;
    use crate::wait::Bound;
    let limit = u64::from(kani::any::<u8>());
    let poll = u64::from(kani::any::<u8>());
    kani::assume(poll >= 1);
    let b = Bound::new(Duration::from_nanos(limit), Duration::from_nanos(poll));
    assert!(b.is_paced());
    let deadline = b.deadline(Instant::ZERO).as_nanos();
    let most = b.max_probes().unwrap();
    assert!(reached(limit, poll, 0, 0));
    let sleeps = u64::from(kani::any::<u16>());
    let now = u64::from(kani::any::<u16>());
    kani::assume(reached(limit, poll, sleeps, now));
    // One probe before each sleep, and the one that did not succeed now.
    let probes = sleeps + 1;
    if now >= deadline {
        assert!(probes < most);
        assert!(now >= limit);
    } else {
        let slept = u64::from(kani::any::<u8>());
        kani::assume(slept >= poll);
        assert!(probes < most);
        assert!(reached(limit, poll, sleeps + 1, now + slept));
    }
}

/// A clock that a wait can show after this many sleeps of at least `poll`:
/// the last one began before the limit.
fn reached(limit: u64, poll: u64, sleeps: u64, now: u64) -> bool {
    now >= sleeps * poll && (sleeps == 0 || (sleeps - 1) * poll < limit)
}

/// `Backoff::next_interval` never shrinks the interval, doubles it only
/// while it is below the cap, and so never takes it past twice the cap
/// unless it started there, for every interval and cap up to 4.29 s (the
/// proptest in `wait` covers the full range).
#[kani::proof]
fn backoff_interval_doubles_up_to_the_cap() {
    use crate::wait::Bound;
    let slept = u64::from(kani::any::<u32>());
    let max = u64::from(kani::any::<u32>());
    let b = Bound::new(Duration::ZERO, Duration::ZERO).backoff(Duration::from_nanos(max));
    let slept = Duration::from_nanos(slept);
    let next = b.next_interval(slept);
    assert!(next >= slept);
    if slept < b.max {
        assert_eq!(next, slept.saturating_mul(2));
        assert!(next < b.max.saturating_mul(2) || next == Duration::MAX);
    } else {
        assert_eq!(next, slept);
    }
}

/// The backoff loop (`wait::Paced`'s: look, stop at the deadline,
/// sleep the interval cut to the deadline, double it) under a clock that
/// advances exactly by each sleep makes its last look exactly at the
/// deadline, and never looks more often than a fixed-interval wait under
/// the same bound would (`max_probes`).
///
/// By induction, as above. The interval is never below `poll`, and never
/// above both `poll` and twice the cap.
#[kani::proof]
fn backoff_loop_lands_on_the_deadline() {
    use crate::wait::{Bound, Pace};
    let limit = u64::from(kani::any::<u8>());
    let poll = u64::from(kani::any::<u8>());
    let max = u64::from(kani::any::<u8>());
    kani::assume(poll >= 1);
    let b = Bound::new(Duration::from_nanos(limit), Duration::from_nanos(poll))
        .backoff(Duration::from_nanos(max));
    let most = b.bound.max_probes().unwrap();
    let valid = |sleeps, now, interval: u64| {
        interval >= poll
            && interval <= poll.max(2 * max)
            && now <= limit
            && (reached(limit, poll, sleeps, now)
                || now == limit && reached(limit, poll, sleeps, sleeps * poll))
    };
    assert!(valid(0, 0, b.bound().poll.as_nanos() as u64));
    let sleeps = u64::from(kani::any::<u16>());
    let now = u64::from(kani::any::<u16>());
    let interval = u64::from(kani::any::<u16>());
    kani::assume(valid(sleeps, now, interval));
    let looks = sleeps + 1;
    assert!(looks <= most);
    if now >= limit {
        assert_eq!(now, limit);
    } else {
        let next = b.next(Duration::from_nanos(interval)).as_nanos() as u64;
        assert!(valid(sleeps + 1, now + interval.min(limit - now), next));
    }
}

/// `DescRing::restore` rebuilds exactly the state a ring reports, for
/// every reachable (head, rung tail, tail) on a small ring, and rejects
/// (leaving the ring unchanged) every triple whose rung tail is not
/// between head and tail.
#[kani::proof]
#[kani::unwind(6)]
fn desc_ring_restore_round_trips() {
    let size: u32 = kani::any();
    kani::assume(size >= 2 && size <= 4);
    let mk = || DescRing::new(HostDma::new([0u8; 4], BusAddr(0)), size, DynShift(0), 1).unwrap();
    let (head, rung, tail): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
    kani::assume(head < 8 && rung < 8 && tail < 8);
    let mut r = mk();
    let ok = r.restore(head, rung, tail);
    let fifo = |a: u32, b: u32| (b + size - a) % size;
    let valid = head < size && rung < size && tail < size && fifo(head, rung) <= fifo(head, tail);
    assert_eq!(ok, valid);
    if ok {
        assert_eq!(
            (r.head().0, r.rung_tail().0, r.tail().0),
            (head, rung, tail)
        );
        assert_eq!(r.needs_doorbell(), rung != tail);
        assert_eq!(r.len(), fifo(head, tail));
        // Reported again, the state restores to itself.
        let mut s = mk();
        assert!(s.restore(r.head().0, r.rung_tail().0, r.tail().0));
        assert_eq!(s.ring(), r.ring());
        assert_eq!(s.rung_tail(), r.rung_tail());
    } else {
        assert!(r.is_empty() && !r.needs_doorbell());
    }
}

/// From any state, a device index releases exactly the words up to the first
/// position with that index, and nothing that was not published.
#[kani::proof]
fn word_ring_release_by_index() {
    let mut r = WordRing::<_, u32>::any(HostDma::new([0u8; 32], BusAddr(0)), 8);
    let (head, rung) = (r.head(), r.published());
    let index: u32 = kani::any();
    if r.release_index(index) {
        assert!(index < 8 && r.head() >= head && r.head() <= rung);
        assert_eq!(r.index(r.head()), index);
        assert!(r.head() - head < 8);
    } else {
        assert_eq!(r.head(), head);
        assert!(index >= 8 || (u64::from(index).wrapping_sub(head) & 7) > rung - head);
    }
}

/// From any state, a batch that is committed adds its words and one that is
/// dropped adds nothing. The state stays one that [`WordRing::any`] knows,
/// which is what lets the proof above start from there.
#[kani::proof]
#[kani::unwind(4)]
fn word_ring_batch_keeps_the_state() {
    let mut r = WordRing::<_, u32>::any(HostDma::new([0u8; 16], BusAddr(0)), 4);
    let (head, rung, tail) = (r.head(), r.published(), r.tail());
    let (asked, pushed): (u32, u32) = (kani::any(), kani::any());
    kani::assume(pushed <= 2);
    let room = r.free();
    let Some(mut b) = r.batch(asked) else {
        assert!(asked > room);
        return;
    };
    for _ in 0..pushed {
        b.push(0);
    }
    let done = if kani::any() { b.commit() } else { None };
    if let Some(end) = done {
        assert!(pushed <= asked);
        assert_eq!(end, tail + u64::from(pushed));
    }
    assert_eq!(r.tail(), done.unwrap_or(tail));
    assert_eq!((r.head(), r.published()), (head, rung));
    assert!(r.tail() - head < 4);
    r.publish(&NopHal::new(), |t| assert_eq!(t, done.unwrap_or(tail)));
    assert_eq!(r.published(), r.tail());
}
