//! Shared DMA intervals and pointer precision.
use super::Pointer;
use crate::{Register, Span};
use hw::BusAddr;

#[kani::proof]
fn split_pointer() {
    let addr: u64 = kani::any();
    let size = usize::from(kani::any::<u16>());
    let shift: u8 = kani::any();
    let split: bool = kani::any();
    let p = Pointer {
        low: Register::dword(0, 0),
        high: split.then(|| Register::dword(0, 4)),
        shift,
    };
    if let Ok(span) = Span::new(BusAddr(addr), size, 0, size)
        && let Ok([lo, hi]) = p.encode(span)
    {
        assert!(shift <= 31);
        assert!(((u64::from(hi) << 32) | u64::from(lo)) << shift == addr);
        if !split {
            assert!(hi == 0);
            let last = addr + (size - 1) as u64;
            assert!((last >> shift) >> 32 == 0);
        }
    }
}

#[kani::proof]
fn symmetric_dma_overlap() {
    let a: u64 = kani::any();
    let b: u64 = kani::any();
    let m = usize::from(kani::any::<u16>());
    let n = usize::from(kani::any::<u16>());
    if let (Ok(left), Ok(right)) = (
        Span::new(BusAddr(a), m, 0, m),
        Span::new(BusAddr(b), n, 0, n),
    ) {
        let same = a <= b + (n - 1) as u64 && b <= a + (m - 1) as u64;
        assert!(left.overlaps(right) == same);
        assert!(right.overlaps(left) == same);
    }
}

#[kani::proof]
fn subranges_stay_in_buffer() {
    let base: usize = kani::any();
    let size: usize = kani::any();
    let offset: usize = kani::any();
    let bytes: usize = kani::any();
    if let Ok(span) = Span::new(BusAddr(0), usize::MAX, base, size) {
        let p = span.position(offset, bytes);
        assert!(p.is_ok() == (bytes != 0 && bytes <= size && offset <= size - bytes));
        if let Ok(start) = p {
            assert!(base <= start && start - base == offset);
            assert!(start + bytes <= base + size);
        }
    }
}
