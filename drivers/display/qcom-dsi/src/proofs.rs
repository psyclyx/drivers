//! Bounds at the host packet boundary.
use crate::wire::{embedded, length, next};
use dsi::Header;

#[kani::proof]
fn header() {
    let h = Header {
        id: kani::any(),
        data: kani::any(),
        long: kani::any(),
    };
    let bta: bool = kani::any();
    let [a, b, c, d] = embedded(h, bta).to_le_bytes();
    assert_eq!([a, b], h.data);
    assert_eq!(c, h.id);
    assert_eq!(d & 0x80, 0x80);
    assert_eq!(d & 0x20 != 0, bta);
    assert_eq!(d & 0x40 != 0, h.long);
}
#[kani::proof]
fn padding() {
    let h = Header {
        id: 0,
        data: kani::any(),
        long: kani::any(),
    };
    let len = length(h);
    assert!(len >= h.payload() + 4 && len < h.payload() + 8 && len % 4 == 0);
}
#[kani::proof]
fn extension() {
    let total = usize::from(kani::any::<u16>());
    let done = usize::from(kani::any::<u16>());
    kani::assume(done < total);
    let n = next(done, total);
    assert!(done < n && n <= total && n - done <= 14);
    if done == 0 {
        assert!(n <= 10);
    }
    let start = n.saturating_sub(14);
    assert!(start <= done && n - start <= 14);
}

#[kani::proof]
fn video_window() {
    let total: u16 = kani::any();
    let porch: u16 = kani::any();
    let offset: u16 = kani::any();
    let line = crate::wire::schedule(total, porch, offset);
    if porch == 0 || porch > total {
        assert!(line.is_err());
        return;
    }
    let word = line.unwrap();
    assert_eq!(word >> 16, 1 << 12);
    let pos = word & 65535;
    assert!(pos > u32::from(total - porch) && pos <= u32::from(total));
    if offset != 0 && offset < porch {
        assert_eq!(pos, u32::from(total - porch) + u32::from(offset));
    } else {
        assert_eq!(pos, u32::from(total - porch) + 1);
    }
}

#[kani::proof]
fn max_return_prefix() {
    let count: u16 = kani::any();
    let id: u8 = kani::any();
    let [lo, hi, kind, flags] = crate::wire::read_prefix(id, count).to_le_bytes();
    assert_eq!(u16::from_le_bytes([lo, hi]), count);
    assert_eq!(kind >> 6, id >> 6);
    assert_eq!(kind & 63, dsi::ty::MAX_RETURN);
    assert_eq!(flags, 0);
}

#[kani::proof]
fn fifo_capacity() {
    use crate::wire::{FIFO_BYTES, can_append};
    let used: usize = kani::any();
    let h = Header {
        id: kani::any(),
        data: kani::any(),
        long: kani::any(),
    };
    let flags = dsi::Flags {
        last: kani::any(),
        lp: kani::any(),
        ack: kani::any(),
    };
    let read: bool = kani::any();
    let lp: bool = kani::any();
    if can_append(used, lp, h, flags, read) {
        assert!(!read && !flags.ack && flags.lp == lp);
        assert!(used + length(h) <= FIFO_BYTES);
        assert!((used + length(h)).next_multiple_of(8) <= FIFO_BYTES);
    } else if flags.lp == lp && !flags.ack && !read {
        assert!(used > FIFO_BYTES || length(h) > FIFO_BYTES - used);
    }
}

#[kani::proof]
fn oscillator_bounds() {
    let f: u32 = kani::any();
    if let Ok(v) = crate::pll::oscillator(f) {
        assert!(v >= 1_000_000_000 - 147 && v <= 3_500_000_000);
        let scaled = u64::from(f) * 38_400_000;
        assert!(u64::from(v) << 18 <= scaled);
        assert!(scaled < (u64::from(v) + 1) << 18);
    }
}
#[kani::proof]
fn divider_bounds() {
    let vco: u32 = kani::any();
    let out: u8 = kani::any();
    let bit: u8 = kani::any();
    let source: u8 = kani::any();
    let pixel: u8 = kani::any();
    if let Ok(r) = crate::pll::Rates::decode(vco, out, bit, source, pixel) {
        assert!(bit > 0 && bit <= 15 && pixel > 0 && pixel <= 15 && source < 4 && out < 4);
        assert!(r.bit <= r.vco >> out);
        assert!(r.byte <= r.bit);
        assert!(r.pixel <= r.vco >> out);
    } else {
        assert!(bit == 0 || bit > 15 || pixel == 0 || pixel > 15 || source >= 4 || out >= 4);
    }
}
