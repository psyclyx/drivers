//! Page entry decoding, aperture and invalidation bounds.
use crate::wire;
#[kani::proof]
fn leaf() {
    let size = match kani::any::<u8>() {
        0 => wire::LARGE,
        1 => wire::SECTION,
        _ => wire::SMALL,
    };
    let mask = size - 1;
    let pa = kani::any::<u64>() & (wire::LIMIT - 1) & !mask;
    let va: u64 = kani::any();
    let attrs = kani::any::<u32>() & 0x7c;
    let pte = wire::leaf(pa, size, attrs);
    assert_eq!(wire::address(pte, size, va), pa | (va & mask));
}
#[kani::proof]
fn invalidate() {
    let first = kani::any::<u64>() & (wire::LIMIT - 1);
    let last = kani::any::<u64>() & (wire::LIMIT - 1);
    let regs = wire::invalidate(first, last);
    assert_eq!(u64::from(regs[0]) << 4, first & !4095);
    assert_eq!(u64::from(regs[1] & !1) << 4, last & !4095);
    assert_eq!(regs[1] & 1, 1);
}
#[kani::proof]
fn cover() {
    let va: u64 = kani::any();
    let pa: u64 = kani::any();
    let len: u64 = kani::any();
    if let Ok((a, b, n)) = wire::cover(va, pa, len) {
        assert_eq!(va - a, pa - b);
        assert!(a + n <= wire::LIMIT && b + n <= wire::LIMIT);
        assert!(n >= len && n - len < 8192 && n != 0);
        assert_eq!((a | b | n) & 4095, 0);
    }
}

#[kani::proof]
fn stream_words() {
    use crate::{Mode, Stream};
    let mode = if kani::any() {
        Mode::System
    } else {
        Mode::Pcie
    };
    let index: u8 = kani::any();
    let pmmu: u8 = kani::any();
    let words: [u32; 4] = kani::any();
    if let Ok(s) = Stream::decode(mode, pmmu, index, words) {
        assert!(s.pmmu < 8 && s.index < 255);
        assert_eq!(s.words(mode).unwrap(), words);
        assert_eq!(words[0] & !0xffff_017f, 0);
        assert_eq!(words[1] & !0x301, 0);
        if mode == Mode::Pcie {
            assert_eq!(words[0] & 256, 0);
            assert_eq!(words[1] & 1, 0);
        }
        if index == 0 {
            assert!(s.filter.is_none());
        }
        assert!(s.tlb.burst.is_power_of_two() && s.tlb.burst <= 64);
    }
}
