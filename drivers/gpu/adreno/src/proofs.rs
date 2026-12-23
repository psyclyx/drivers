//! Bounded proofs.
use crate::chip::Span;
use crate::pm4;
use crate::regs::CpProtect;

/// Header parity makes each half-field odd, for every opcode and count.
#[kani::proof]
fn type7_headers_have_odd_parity() {
    let h = pm4::type7(kani::any(), kani::any());
    assert!(h >> 28 == 7);
    assert!((h >> 16 & 0xff).count_ones() % 2 == 1);
    assert!((h & 0xffff & !(1 << 14)).count_ones() % 2 == 1);
    assert!(h & (1 << 14 | 0xf << 24) == 0);
}

/// The same for register writes. The register number survives.
#[kani::proof]
fn type4_headers_have_odd_parity() {
    let reg: u32 = kani::any();
    kani::assume(reg < 1 << 18);
    let h = pm4::type4(reg, kani::any());
    assert!(h >> 28 == 4);
    assert!((h >> 8 & 0xf_ffff).count_ones() % 2 == 1);
    assert!((h & 0xff).count_ones() % 2 == 1);
    assert!(h >> 8 & 0x3_ffff == reg);
}

/// No length can set the bit that makes a stream privileged.
#[kani::proof]
fn a_stream_is_never_privileged() {
    let packet = pm4::indirect_buffer(kani::any(), kani::any());
    assert!(packet[3] >> 20 == 0);
}

/// A span either encodes exactly or not at all.
#[kani::proof]
fn protection_spans_encode_exactly() {
    let span = Span {
        first: kani::any(),
        last: kani::any(),
        secret: kani::any(),
    };
    if let Some(p) = span.encode() {
        assert!(p.get(CpProtect::BASE_ADDR) == span.first);
        assert!(span.first + p.get(CpProtect::MASK_LEN) == span.last);
        assert!(p.is_set(CpProtect::READ) == span.secret);
    } else {
        assert!(span.last > 0x3_ffff || span.last < span.first || span.last - span.first > 0x1fff);
    }
}

/// Only the three fused values select anything, and never a level faster
/// than the bin's.
#[kani::proof]
#[kani::unwind(5)]
fn speed_bins_select_or_refuse() {
    use crate::{Chip, ChipId, Variant};
    let chip = Chip::find(ChipId(0x0601_0900), Variant::Wrapper).unwrap();
    let fuse: u8 = kani::any();
    match chip.levels(fuse) {
        Ok(levels) => {
            let top = levels[0].hz;
            assert!(fuse != 0 || top == 875_000_000);
            assert!(fuse != 138 || top == 650_000_000);
            assert!(fuse != 92 || top == 430_000_000);
            assert!(fuse == 0 || fuse == 138 || fuse == 92);
        }
        Err(_) => assert!(fuse != 0 && fuse != 138 && fuse != 92),
    }
}

/// `N` full submissions and the boot packets leave a word free.
#[kani::proof]
fn full_queue_fits_the_ring() {
    let (n, s): (usize, usize) = (kani::any(), kani::any());
    kani::assume(n <= 1024 && s < 256);
    // The queue's own condition.
    kani::assume(n * crate::words(s) + 64 < crate::RING_WORDS as usize);
    let used = 32 + n * crate::words(s);
    assert!(used <= crate::RING_WORDS as usize - 1);
}
