//! Kani bounded proofs for the pure building blocks.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`). Each harness states a
//! property over *all* inputs of the given bit width, so where a proptest
//! samples, these exhaust.

#![allow(dead_code)]

use crate::array_mmio::ArrayMmio;
use crate::bits::{Bits, Field, Register};
use crate::dma::{BusAddr, HostDma, Segment};
use crate::hal::NopHal;
use crate::mmio::Reg;
use crate::ring::{DescRing, DynShift, PhaseRing, Ring, Slot};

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
/// for every small geometry and every reachable claim count.
#[kani::proof]
#[kani::unwind(6)]
fn desc_ring_offsets_and_doorbell() {
    let size: u32 = kani::any();
    kani::assume(size >= 2 && size <= 4);
    let shift: u8 = kani::any();
    kani::assume(shift <= 2);
    // 4 entries of at most 4 bytes.
    let mut r = DescRing::new(
        HostDma::new([0u8; 16], BusAddr(0x100)),
        size,
        DynShift(shift),
        1,
    )
    .unwrap();
    let hal = NopHal::<ArrayMmio<1>, HostDma<[u8; 16]>>::new();
    let mmio = ArrayMmio::<1>::new();
    let db = Reg::<u32>::new(0);
    let n: u32 = kani::any();
    kani::assume(n <= 4);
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
