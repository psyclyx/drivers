use crate::wire;
#[kani::proof]
fn colors() {
    let exponent: u32 = kani::any();
    kani::assume(exponent > 0 && exponent <= 15);
    let n = 1u32 << exponent;
    let (head, tail, device): (u16, u16, u16) = kani::any();
    if let Some(done) = wire::completed(n, head, tail, device) {
        assert!(u32::from(head) < n * 2 && u32::from(tail) < n * 2 && u32::from(device) < n * 2);
        assert!(done < n);
        assert_eq!((u32::from(head) + done) % (2 * n), u32::from(device));
    }
}

#[kani::proof]
fn encoded_block() {
    let v: u64 = kani::any();
    if let Some(s) = wire::block(v) {
        assert!(s.len.is_power_of_two() && s.len >= 64 && s.len <= 4096);
        assert!(s.addr.is_aligned(u64::from(s.len)));
        assert_eq!(wire::encode_block(s), Some(v));
    }
}
#[kani::proof]
fn region() {
    let a = hw::BusAddr(kani::any());
    let n: u64 = kani::any();
    if wire::address(a, n) {
        assert!(n > 0 && a.0 + n <= wire::LIMIT);
    }
}
#[kani::proof]
fn descriptor() {
    let split: bool = kani::any();
    let layout = if split {
        wire::Layout::Split
    } else {
        wire::Layout::Page
    };
    let word: u64 = kani::any();
    if let Ok(o) = layout.decode(word, kani::any()) {
        assert!(o.offset() + o.bytes() <= if split { 3072 } else { 4096 });
        if let wire::Outcome::Compressed { bytes, hash, .. } = o {
            assert!(bytes > 0);
            assert_eq!(bytes, (word >> 16) as u16);
            assert_eq!(hash, (word >> 32) as u32);
        }
    }
}
#[kani::proof]
fn source_block() {
    let s = hw::Segment::new(hw::BusAddr(kani::any()), kani::any());
    if let Some(v) = wire::source(s) {
        assert!((1..=7).contains(&(v >> 60)));
        let size = 32u64 << (v >> 60);
        assert!(size >= u64::from(s.len) && s.len > 0);
        assert!(size <= wire::PAGE as u64 && s.addr.is_aligned(size));
        assert_eq!(s.addr.0, v & 0x00ff_ffff_ffff);
    }
}
